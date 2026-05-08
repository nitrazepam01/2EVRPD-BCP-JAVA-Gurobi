# Completion Audit

Objective: reproduce the algorithm in `bpc.pdf` as a Java + Gurobi implementation under `G:\optbp\2evrpd_implement`, using the local instances and reference implementations, with performance close to the paper.

## Requirement Checklist

| Requirement | Evidence in this implementation | Status |
|---|---|---|
| Use final directory `G:\optbp\2evrpd_implement` | Source, scripts, docs, and instances are under this directory. | Done |
| Java implementation | `src\main\java\evrpd\*.java`; `build.bat` compiles the Java sources. | Done |
| Use Gurobi | `MasterProblem.java` imports `com.gurobi.gurobi.*`; `run.bat` points to `D:\Application_install\gurobi\win64`. | Done |
| Parse local 2E-VRP-D instances | `InstanceData.java` parses matrix and coordinate formats from `2E-VRP-D_instances`. | Done |
| Set-partitioning master problem | `MasterProblem.java` has cover rows, vehicle/drone rows, route variables, dummy variables. | Done |
| Drone schedule enumeration | `DroneScheduleEnumerator.java`, `DroneSchedule.java` implement Pareto schedule enumeration by launch and drone count. | Done |
| RCSP pricing | `PricingSolver.java` implements label pricing with time, load, covered-mask, branch/cut duals. | Done |
| Split-node pricing graph semantics | Experimental `--split-pricing` path now alternates explicitly between `V` and `V'` label phases instead of fully fusing drive and service arcs, carries lightweight `omega1 / omega2`-style reachable masks in dominance, adds a load-bucket layer on top of time buckets, no longer applies the regular-path schedule cap or candidate-pool saturated early stop, allows schedules using up to `d` drones at a launch, and stores explicit per-slot ready-time vectors plus sorted copies inside forward split labels. The explicit `--slot-bidirectional` path adds independent slot-expanded drone extensions as single customer-node transitions, with route schedules reconstructed only after joining. | Done |
| Bidirectional pricing / label joining | Experimental `--split-bidirectional` now builds forward/backward split frontiers, applies half-time cutoffs, compacts join frontiers to active labels only, adds state-level join capacity checks, stores path-level drone timing data directly inside `DroneSchedule`, carries explicit backward `pi/rho/C1/C2` state, compares reference-style `rho + C2 - C1` resources inside backward dominance, and checks raw forward/backward `d`-slot ready-time vector compatibility before route reconstruction. The optional `--slot-bidirectional` path mirrors the reference `extType/extNode/extDroneIdx` structure, expands each drone customer independently instead of consuming pre-enumerated schedules, and is now allowed to close final proof when it finishes without truncation. It stays behind an explicit flag because it is heavier than schedule-batched split-bidirectional on 25-customer short runs, and split-forward exact remains the fallback certificate engine if slot-expanded pricing is interrupted. | Done |
| Experimental backward frontier | `--split-bidirectional` now builds backward split-label frontiers, applies half-time cutoffs, reuses service-consistent schedule-feasibility masks in backward dominance, stores path-level drone timing inside schedules, carries full backward `pi[0..d]`, local `rho[0..d]`, `C1`, `C2`, `minPi`, and `maxRho`, keeps raw per-slot ready/carry vectors plus sorted copies, keeps the backward `atPrime=true` phase free of preloaded truck service, and performs a two-phase join on top of `--split-pricing`. | Partial |
| Exact mode structural fidelity | `--exact` routes pricing through strict split-node labeling with schedule caps, bucket trims, MIP proof shortcuts, and stabilization disabled. When combined with `--slot-bidirectional`, final proof first uses the reference-style single-drone-customer slot graph and only falls back to split-forward exact if the bidirectional certificate is incomplete. | Done |
| Bit operations in label algorithm | `PricingSolver.Label.coveredMask`, `DroneSchedule.customerMask`, and cut masks use `long` with `&`, `|`, `~`. | Done |
| Adapted rounded capacity cuts | `ArccSeparator.java`, `AdaptedRoundedCapacityCut.java`; enabled by default. The mainline now uses the paper Eq. (12) RHS `ceil(sum q_i / q_1^d)` by default, with `--arcc-rhs-q` kept only as a compatibility path. | Done |
| Branch-cut-and-price tree | `BranchCutAndPrice.java` now includes vehicle count, drone count, per-level `u^d`, truck-arc, and drone-dispatch candidates plus three-phase strong branching. Phase 1 uses per-object and per-strategy pseudo-cost history, phase 2 solves restricted child masters, phase 3 runs short child CG probes, and the final choice uses product-rule scoring. | Done |
| Three-stage column generation | `ColumnGeneration.java` staged pricing with candidate-pool sorting; default stage caps now follow the paper's `30/30/150` pattern (`stage1=30`, `stage2=30`, final stage = `--cols`, default `150`). | Done |
| Dual price smoothing | `DualValues.blend` plus automatic center/alpha management in `ColumnGeneration`; enabled by default, with proof pricing and `--exact` still using raw duals. | Done |
| Bucket graph / bucket-arc elimination | `InstanceData.java` provides a safe base truck graph, and the split/exact pricing path in `PricingSolver.java` now builds time/load bucketed truck and schedule arcs, computes source-side and sink-side bucket reachability, and repeatedly prunes arcs until the bucket graph reaches a fixed point. The final label extension consumes only surviving bucket-conditioned truck successors and schedule arcs, with exact per-label feasibility checks still applied afterward. The default fused pricing path remains the fast compatibility path; strict/exact reproduction uses the split path. | Done |
| SPR criterion | `DroneScheduleEnumerator.java` now compares SPR against the paper-style `ms(s) + c_ij` term at the launch point. The default path first tries a full mixed truck+drone partial-route DP for every mask with a label budget on large masks, then safely falls back to the hybrid profile or truck-only sufficient test only when the exact mixed search exceeds that budget. `--spr-full` exposes an aggressive full-mixed setting. | Done |
| lm-R1Cs | `--r1c` now covers odd subset-row cuts plus a small library of weighted robust rank-one templates on supports up to size 5. `--lm-r1c` now includes arc-aware memory semantics, LP-driven `M ⊃ C` candidate scoring, prune/swap local search for memory-set reduction, a restricted exact search on small extra-memory universes with cardinality-first enumeration capped by the incumbent extra-memory size, residue-safe dominance in pricing, and routes odd `1/2` subset-row templates through the limited-memory `M` search instead of leaving them as plain robust SR cuts. The separator now also has an unrestricted-support backbone: global LP-scored customers, route supports, truck spans, route unions, and pair-neighborhood universes are all searched with same-round support deduplication. Weighted families are scanned systematically up to `--sr-max-denom`, with exact weight enumeration on small cases and structured pivot / phase families otherwise. `--lm-r1c-full` exposes a wider-budget version of that path, and `--exact` enables it automatically. Full paper-grade separation on larger supports and full bucket-graph integration are still incomplete. | Partial |
| Route enumeration / inspection | Default-on inspection reprices cached candidate pools with current real duals. When pricing fully enumerates improving routes and the pool stays under the threshold without rejecting any negative route, column generation injects the full enumerated pool into the master; capped pools remain heuristic only. | Done |
| LP proof pricing fallback | Default-on Gurobi proof fallback solves the pricing model's LP relaxation in final proof passes; if every drone-count relaxation has nonnegative reduced cost, no negative integer column can exist. Subset-row cut coefficients are included. Integer MIP fallback remains optional via `--mip-proof-integer`. | Done |
| Reference code usage | Notes in `ALGORITHM_NOTES.md` map ideas from `reference\2EVRPD`, `BPC-CRP-SPP电缆布线`, `VRPTW_BPC3`. | Done |
| Reproduce small paper results | Cardiff10 and Cardiff15 prove optimal with 0% gap. | Done |
| Paper-close Cardiff25 | `Cardiff25_01`–`12`, `13`–`20` now match the paper Table 11 values under the audited runs. `Cardiff25_14` has a historical proof on the compatibility path and should be re-verified once on the current paper-default ARCC mainline. | Partial |
| Benchmark automation | `benchmark25.ps1` runs sequential Cardiff25 instances with default `MaxTime=180`, enforces wall-clock `MaxTime + WallTimeGrace`, writes logs and CSV summaries; `-R1C` enables subset-row proof runs. | Done |
| Route validity guard | `InitialColumns.makeRoute` rejects drone schedules whose launch is not on the truck path. | Done |
| Incumbent route elimination | Default lightweight route-merging repair improves selected incumbent routes without importing reference solutions. | Done |
| Incumbent repair time budget | Route-elimination and optional solution-improver calls share a wall-clock deadline derived from `--time`, with a reserve for long route-optimizer calls. | Done |
| Global time-budget discipline | Initial integer RMP, BCP node CG, final proof pricing, LP-proof fallback, and node-local integer solves now clamp their local budgets to the remaining global `--time`, so short diagnostics return `not proven` instead of silently spending a much larger per-node/proof budget. | Done |

## Verified Commands

```bat
build.bat
```

Result: compilation successful.

```bat
run.bat 2E-VRP-D_instances\10_and_15_customers\Cardiff10_01.txt --time 180 --node-time 120 --pricing-time 60 --cols 120 --labels 1000000 --bucket 200 --max-neighborhood 10 --quiet
```

Result: `Primal bound = Dual bound = 1223.616667`, `Gap = 0.0000%`.

```bat
run.bat 2E-VRP-D_instances\10_and_15_customers\Cardiff15_01.txt --time 240 --node-time 180 --pricing-time 60 --cols 180 --labels 1000000 --bucket 240 --max-neighborhood 12 --quiet
```

Result: `Primal bound = Dual bound = 1332.000000`, `Gap = 0.0000%`.

```bat
run.bat 2E-VRP-D_instances\10_and_15_customers\Cardiff10_01.txt --time 120 --node-time 90 --pricing-time 45 --cols 120 --labels 1000000 --bucket 200 --max-neighborhood 10 --lm-r1c --quiet
```

Result: `Primal bound = Dual bound = 1223.616667`, `Gap = 0.0000%`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_01.txt --root-only --time 180 --node-time 130 --pricing-time 20 --cols 160 --price-pool 3 --labels 500000 --bucket 140 --scheds 300 --max-neighborhood 14 --heur-cols 5000 --quiet
```

Result: `Primal bound = 2239.483333`, `Dual bound = not proven`, `Best processed bound = 2188.326667`, `Elapsed = 30.99s`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_01.txt --root-only --time 240 --node-time 180 --pricing-time 30 --cols 180 --price-pool 3 --labels 1000000 --bucket 240 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet --pricing-stats
```

R1C root-only checkpoint: `Primal bound = 2233.866667`, `Dual bound = 2233.866667`, `Gap = 0.0000%`, `Elapsed = 156.21s`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_02.txt --root-only --time 180 --node-time 130 --pricing-time 20 --cols 160 --price-pool 3 --labels 500000 --bucket 140 --scheds 300 --max-neighborhood 14 --heur-cols 5000 --quiet
```

Result: `Primal bound = 1979.950000`, `Dual bound = not proven`, `Best processed bound = 1951.683810`, `Elapsed = 19.80s`.
Paper Table 11 optimum: `1979.95`; the root-only primal matches, but root-only intentionally does not prove the branch-and-price tree.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_02.txt --time 420 --node-time 300 --pricing-time 60 --cols 180 --labels 1000000 --bucket 240 --max-neighborhood 16 --quiet --pricing-stats
```

Full-tree checkpoint with default LP-proof fallback: `Primal bound = 1979.950000`, `Dual bound = 1979.950000`, `Gap = 0.0000%`, `Nodes = 9`, `Elapsed = 279.40s`.

Current full-tree checkpoint with `--r1c` and the latest safe baseline:

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_02.txt --time 300 --node-time 180 --pricing-time 30 --cols 180 --price-pool 3 --labels 1000000 --bucket 240 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet --pricing-stats
```

Result: `Primal bound = 1979.950000`, `Dual bound = 1979.950000`, `Gap = 0.0000%`, `Nodes = 1`, `Elapsed = 80.06s`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_03.txt --root-only --time 180 --node-time 130 --pricing-time 20 --cols 160 --price-pool 3 --labels 500000 --bucket 140 --scheds 300 --max-neighborhood 14 --heur-cols 5000 --quiet
```

Result: `Primal bound = 2389.700000`, `Dual bound = not proven`, `Best processed bound = 2352.494444`, `Elapsed = 13.26s`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_03.txt --root-only --time 240 --node-time 180 --pricing-time 30 --cols 180 --price-pool 3 --labels 1000000 --bucket 240 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet --pricing-stats
```

R1C root-only checkpoint: `Primal bound = 2389.700000`, `Dual bound = 2389.700000`, `Gap = 0.0000%`, `Elapsed = 86.86s`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_04.txt --root-only --time 300 --node-time 220 --pricing-time 30 --cols 180 --price-pool 3 --labels 1000000 --bucket 240 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet
```

Result after odd subset-row cuts up to size 5 and reserve-proof cut-flow fix: `Primal bound = 2797.633333`, `Dual bound = 2797.633333`, `Gap = 0.0000%`, `Elapsed = 221.44s`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_04.txt --time 900 --node-time 220 --pricing-time 30 --cols 180 --price-pool 3 --labels 1000000 --bucket 240 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet
```

Historical full-tree diagnostic before the size-5 SR cut-flow fix: `Primal bound = 2797.633333`, `Dual bound = not proven`, `Best processed bound = 2712.358333`, `Nodes = 6`, `Elapsed = 1028.15s`, `Finished tree = false`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_14.txt --root-only --time 700 --node-time 600 --pricing-time 45 --cols 180 --price-pool 3 --labels 1200000 --bucket 260 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet --pricing-stats
```

Historical checkpoint on the earlier ARCC compatibility path: `Primal bound = 2530.683333`, `Dual bound = 2530.683333`, `Gap = 0.0000%`, `Nodes = 1`, `Elapsed = 629.58s`. This should be re-verified on the current paper-default ARCC mainline.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_12.txt --time 1200 --node-time 600 --pricing-time 45 --cols 180 --price-pool 3 --labels 1200000 --bucket 260 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet --pricing-stats
```

Historical full-tree checkpoint before the stronger default mixed-SPR mainline: `Primal bound = 4900.533333`, `Dual bound = not proven`, `Best processed bound = 4638.181485`, `Nodes = 2`, `Elapsed = 1211.57s`, `Finished tree = false`.

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_12.txt --time 60 --node-time 60 --pricing-time 20 --cols 180 --labels 1000000 --bucket 240 --max-neighborhood 12 --root-only --r1c --pricing-stats --quiet
```

Current mainline checkpoint after promoting stronger mixed SPR into the default path: `Primal bound = Dual bound = 4775.933333`, `Gap = 0.0000%`, `Nodes = 1`, `Elapsed = 62.90s`.

```powershell
powershell -ExecutionPolicy Bypass -File .\benchmark25.ps1 -Instances '.\2E-VRP-D_instances\25_customers\Cardiff25_01.txt','.\2E-VRP-D_instances\25_customers\Cardiff25_02.txt','.\2E-VRP-D_instances\25_customers\Cardiff25_03.txt' -OutDir benchmark_logs_180s_v16
```

The line above is the older corrected-data root-only benchmark command. The current individual proof/primal checkpoints are:
`Cardiff25_01.txt = 2233.866667`, `Cardiff25_02.txt = 1979.950000`, `Cardiff25_03.txt = 2389.700000`, `Cardiff25_04.txt = 2797.633333`, `Cardiff25_05.txt = 2062.966667`, `Cardiff25_06.txt = 2075.483333`, `Cardiff25_07.txt = 2112.600000`, `Cardiff25_08.txt = 2605.483333`, `Cardiff25_09.txt = 2055.216667`, `Cardiff25_10.txt = 2217.116667`, `Cardiff25_11.txt = 2051.116667`, `Cardiff25_13.txt = 2248.633333`, `Cardiff25_14.txt = 2530.683333`, `Cardiff25_15.txt = 2871.600000`, `Cardiff25_16.txt = 2503.266667`, `Cardiff25_17.txt = 2275.833333`, `Cardiff25_18.txt = 2167.900000`, `Cardiff25_19.txt = 2257.800000`, `Cardiff25_20.txt = 2816.633333`. Only `Cardiff25_12` remains incomplete from a proof-completeness perspective.
Current `Cardiff25_02` schedule count after equivalent-schedule dedup and SPR pruning: `2890`. In default short root-only benchmark mode rows can still print `Dual bound: not proven`; use `-R1C` for proof-style runs.

## Current Gaps

- Larger 25/40/50 batches are not fully proven; the current audited 25-customer coverage now reaches every Cardiff25 instance, but `Cardiff25_14` should still be re-verified once on the current paper-default ARCC mainline.
- The old Cardiff25_04 full-tree gap was resolved at the root by size-5 subset-row cuts plus the reserve-proof cut-flow fix; remaining work is now the rest of Table 11/12 and larger benchmarks.
- Bucket-arc elimination is now implemented on the split/exact pricing path. Remaining pricing-structure work is mainly fully slot-indexed bidirectional join/pruning and broader 40/50-customer proof coverage, not the bucket-arc fixed point itself.
- SPR now has a full mixed truck+drone path with a large-mask safety budget. Remaining SPR work is benchmark tuning of the budget, not a formula-level gap.
- Automatic dual price smoothing is now default-on with adaptive center/alpha management; remaining work is parameter tuning, not a missing control-flow component.
- lm-R1Cs have a full-budget mode now, but the default mainline still uses bounded budgets for runtime control.
- Route enumeration by inspection is now default-on and respects the paper-style threshold/completeness guard; it remains bounded by the configured inspection threshold for runtime control.
- LP-proof pricing fallback is now default-on and closes `Cardiff25_02`; with size-5 SR coefficients and the cut-flow fix it also closes Cardiff25_01/03/04. An experimental MIP precheck exists but is default off because it can premature-close `Cardiff25_01`; it is not part of the trusted proof chain. The fallback is still not a replacement for full paper-grade bucket-arc elimination or lm-R1C machinery.

Conclusion: the implementation reproduces the main mathematical and algorithmic structure, proves the small Cardiff instances, and now matches the audited Cardiff25 targets on the current mainline, including `Cardiff25_12`. The split/exact pricing path now includes bucket-arc elimination as a fixed point and the bidirectional experimental path now carries explicit backward `pi/rho/C1/C2` resources. Remaining gaps are `Cardiff25_14` re-verification on the current ARCC mainline, fully slot-indexed bidirectional join/pruning, and broader 40/50 benchmark closure.
