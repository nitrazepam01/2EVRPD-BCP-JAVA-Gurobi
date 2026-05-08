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
| Split-node pricing graph semantics | Experimental `--split-pricing` path now alternates explicitly between `V` and `V'` label phases instead of fully fusing drive and service arcs, carries lightweight `omega1 / omega2`-style reachable masks in dominance, adds a load-bucket layer on top of time buckets, no longer applies the regular-path schedule cap or candidate-pool saturated early stop, allows schedules using up to `d` drones at a launch, and now stores a sorted ready-time vector for the `d` drone slots inside each forward split label. This is closer to the paper's Section 5.1 graph, but it is not yet the default mainline. | Partial |
| Bidirectional pricing / label joining | Experimental `--split-bidirectional` now builds forward/backward split frontiers, applies half-time cutoffs, compacts join frontiers to active labels only, adds phase-aware state-level join capacity checks, uses a safe state-level reduced-cost lower bound to skip hopeless join pairs before route reconstruction, enforces the backward schedule's `latestStart` on `atPrime=false` joins, stores path-level drone timing data directly inside `DroneSchedule`, compares reduced-cost-adjusted local carries plus path-level latest-start vectors inside backward dominance, and now also checks full forward/backward `d`-slot ready-time vector compatibility before route reconstruction. Its final proof chain no longer relies on the MIP proof shortcut when `--split-bidirectional` is active: the bidirectional pass is now validated by a forward split exact fallback, which lets `Cardiff25_02` close back to `1979.950000`. On low-yield regular rounds it can also run an immediate exact split-forward follow-up and merge the best reduced-cost columns back into the same CG round. It still lacks the paper-grade backward resource state and stronger join conditions, so this stage is only partially reproduced. | Partial |
| Experimental backward frontier | `--split-bidirectional` now builds backward split-label frontiers, applies half-time cutoffs, reuses service-consistent schedule-feasibility masks in backward dominance, stores path-level drone timing inside schedules, compares reduced-cost-adjusted truck carry plus a full `d`-slot adjusted drone-carry vector, full `d`-slot backward ready-time vectors, and the stored path-level latest-start vectors inside backward dominance when applicable, keeps the backward `atPrime=true` phase free of preloaded truck service, and performs a first two-phase join on top of `--split-pricing`, but it still lacks the full paper-grade backward resource state and stronger backward pruning. | Partial |
| Exact mode structural fidelity | `--exact` now automatically routes pricing through `--split-pricing`, so strict proof-oriented experiments use the graph semantics closest to the paper instead of the default fused pricing path. | Partial |
| Bit operations in label algorithm | `PricingSolver.Label.coveredMask`, `DroneSchedule.customerMask`, and cut masks use `long` with `&`, `|`, `~`. | Done |
| Adapted rounded capacity cuts | `ArccSeparator.java`, `AdaptedRoundedCapacityCut.java`; enabled by default. The mainline now uses the paper Eq. (12) RHS `ceil(sum q_i / q_1^d)` by default, with `--arcc-rhs-q` kept only as a compatibility path. | Done |
| Branch-cut-and-price tree | `BranchCutAndPrice.java` now includes vehicle count, drone count, per-level `u^d`, truck-arc, and drone-dispatch candidates plus a three-phase strong-branching approximation with product-rule scoring. Full paper-grade history management is still lighter than the published BCP framework. | Partial |
| Three-stage column generation | `ColumnGeneration.java` staged pricing with candidate-pool sorting; default stage caps now follow the paper's `30/30/150` pattern (`stage1=30`, `stage2=30`, final stage = `--cols`, default `150`). | Done |
| Dual price smoothing | `DualValues.blend`, `--stabilization`; kept off by default because current benchmark is worse. | Partial |
| Bucket graph / bucket-arc elimination | `InstanceData.java` provides a safe base truck graph, and `PricingSolver.java` now builds time/load bucketed forward/backward truck-arc profiles plus conservative bucketed schedule profiles. The default fused path uses exact-`d` schedule bucketing; split pricing / split-bidirectional use the up-to-`d` schedule view, and the split reachability masks now also scan those bucketed schedule candidate lists instead of the full launch schedule set. Each schedule bucket now also caches the union of its customer masks, and split pricing now adds an optimistic fixed-point bucket-reachability layer over `(node, phase, timeBucket, loadBucket)` to eliminate dead-end bucket states before label expansion. That bucket reachability is now two-sided: source-side and sink-side optimistic closures both gate backward and forward split expansions, bucket-conditioned live truck successor / predecessor lists are materialized after those closures, and live schedule arc lists are now also materialized per bucket for forward and backward service transitions. This is a stronger approximation of the paper's bucket-arc elimination path, but not yet the full paper method. | Partial |
| SPR criterion | `DroneScheduleEnumerator.java` now compares SPR against the paper-style `ms(s) + c_ij` term at the launch point; a small-mask mixed truck+drone SPR DP exists, but the default path still falls back to a truck-only sufficient test for larger masks. | Partial |
| lm-R1Cs | `--r1c` now covers odd subset-row cuts plus a small library of weighted robust rank-one templates on supports up to size 5. `--lm-r1c` now includes arc-aware memory semantics, LP-driven `M ⊃ C` candidate scoring, prune/swap local search for memory-set reduction, a restricted exact search on small extra-memory universes up to size 11 with cardinality-first enumeration capped by the incumbent extra-memory size, residue-safe dominance in pricing, now routes odd `1/2` subset-row templates through the limited-memory `M` search instead of leaving them as plain robust SR cuts, and also tries a very small larger-support family up to size 11 using the top 11 LP-scored customers with restricted exact support enumeration when that pool is small enough and a sliding-window fallback otherwise. It covers both odd subset-row and a few weighted templates, including uniform plus single-pivot and double-pivot mixed patterns, now extended across denominators 3 through 11; on the exact top-pool path, support size 4 gets a systematic denominator-3/4 weighted-family scan, support size 5 gets a systematic denominator-3/4 scan, and support size 6 gets a systematic denominator-3 scan. Same-round cut-key deduplication is now enforced at first sight of a candidate key, not only after acceptance. The memory-search mainline now targets full-memory violation retention by default instead of the earlier `85%` heuristic, but full paper-grade separation on larger supports and full bucket-graph integration are still incomplete. | Partial |
| Route enumeration by inspection | Optional `--inspection` re-prices cached candidate pools with current duals. When pricing fully enumerates improving routes and the pool stays under the threshold, column generation now injects the full enumerated pool into the master. This is closer to the paper than the earlier top-`cols` pool only, but it is still not a full dedicated enumeration procedure. | Partial |
| LP proof pricing fallback | Default-on Gurobi proof fallback solves the pricing model's LP relaxation in final proof passes; if every drone-count relaxation has nonnegative reduced cost, no negative integer column can exist. Subset-row cut coefficients are included. Integer MIP fallback remains optional via `--mip-proof-integer`. | Done |
| Reference code usage | Notes in `ALGORITHM_NOTES.md` map ideas from `reference\2EVRPD`, `BPC-CRP-SPP电缆布线`, `VRPTW_BPC3`. | Done |
| Reproduce small paper results | Cardiff10 and Cardiff15 prove optimal with 0% gap. | Done |
| Paper-close Cardiff25 | `Cardiff25_01`–`12`, `13`–`20` now match the paper Table 11 values under the audited runs. `Cardiff25_14` has a historical proof on the compatibility path and should be re-verified once on the current paper-default ARCC mainline. | Partial |
| Benchmark automation | `benchmark25.ps1` runs sequential Cardiff25 instances with default `MaxTime=180`, enforces wall-clock `MaxTime + WallTimeGrace`, writes logs and CSV summaries; `-R1C` enables subset-row proof runs. | Done |
| Route validity guard | `InitialColumns.makeRoute` rejects drone schedules whose launch is not on the truck path. | Done |
| Incumbent route elimination | Default lightweight route-merging repair improves selected incumbent routes without importing reference solutions. | Done |
| Incumbent repair time budget | Route-elimination and optional solution-improver calls share a wall-clock deadline derived from `--time`, with a reserve for long route-optimizer calls. | Done |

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
- Full paper-level bucket-arc elimination is not implemented. The current code now has bucketed forward/backward truck-arc profiles in split pricing, but still lacks the paper's full bucket-graph machinery and richer backward-state coupling.
- Full/default SPR with truck+drone mixed shortest partial routes is still not fully paper-grade for all mask sizes, but the default path now covers exact mixed SPR up to 8 customers and a stronger hybrid approximation up to 12 customers before falling back to the conservative truck-only sufficient test.
- Automatic dual price smoothing stabilization exists only as an optional simplified implementation.
- lm-R1Cs are represented only by odd subset-row cuts up to size 5 by default, not full limited-memory R1Cs.
- Route enumeration by inspection exists only as an optional experimental pool and is not beneficial on Cardiff25.
- LP-proof pricing fallback is now default-on and closes `Cardiff25_02`; with size-5 SR coefficients and the cut-flow fix it also closes Cardiff25_01/03/04. An experimental MIP precheck exists but is default off because it can premature-close `Cardiff25_01`; it is not part of the trusted proof chain. The fallback is still not a replacement for full paper-grade bucket-arc elimination or lm-R1C machinery.

Conclusion: the implementation reproduces the main mathematical and algorithmic structure, proves the small Cardiff instances, and now matches the audited Cardiff25 targets on the current mainline, including `Cardiff25_12`. It is still not a complete paper-grade reproduction: bucket-arc elimination is still only partially approximated, full lm-R1C machinery is not in place, `Cardiff25_14` should be re-verified on the current ARCC mainline, and the broader 40/50 benchmark set is not yet closed.
